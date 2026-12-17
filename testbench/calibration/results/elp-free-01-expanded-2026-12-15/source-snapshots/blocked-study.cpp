// Offline calibration experiments: no camera access or live calibration writes.
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>
using json=nlohmann::json;
namespace fs=std::filesystem;
struct View {std::string id,split,zone,depth;std::vector<cv::Point2f> corners;};
json read(const fs::path& path){std::ifstream s(path);if(!s)throw std::runtime_error("Cannot read "+path.string());json j;s>>j;return j;}
void write(const fs::path& p,const json& j){std::ofstream f(p);if(!f)throw std::runtime_error("Cannot write "+p.string());f<<j.dump(2)<<'\n';}
std::vector<cv::Point3f> board(int cols,int rows,double square){std::vector<cv::Point3f> out;for(int y=0;y<rows;y++)for(int x=0;x<cols;x++)out.emplace_back(x*square,y*square,0);return out;}
json matrix(const cv::Mat& input){cv::Mat m;input.convertTo(m,CV_64F);json out=json::array();for(int y=0;y<m.rows;y++){json row=json::array();for(int x=0;x<m.cols;x++)row.push_back(m.at<double>(y,x));out.push_back(row);}return out;}
json stats(std::vector<double> x){if(x.empty())return nullptr;std::sort(x.begin(),x.end());double sum=std::accumulate(x.begin(),x.end(),0.),s2=0;for(double v:x)s2+=v*v;return {{"n",x.size()},{"mean",sum/x.size()},{"rms",std::sqrt(s2/x.size())},{"p95",x[std::max<size_t>(1,std::ceil(.95*x.size()))-1]},{"max",x.back()}};}
json inspect_image(const cv::Mat& gray,int cols,int rows,double min_spacing){
 if(gray.empty())throw std::runtime_error("PNG decoding failed");
 std::vector<cv::Point2f> points;bool found=cv::findChessboardCornersSB(gray,{cols,rows},points,cv::CALIB_CB_NORMALIZE_IMAGE|cv::CALIB_CB_EXHAUSTIVE|cv::CALIB_CB_ACCURACY);
 json out={{"opencv_version",CV_VERSION},{"found",found},{"accepted",false},{"width",gray.cols},{"height",gray.rows},{"detector","findChessboardCornersSB: NORMALIZE_IMAGE|EXHAUSTIVE|ACCURACY"},{"corners",json::array()}};
 if(!found){out["reason"]="checkerboard_not_detected";return out;}
 std::vector<double> spacings;cv::Point2d centre(0,0);
 for(size_t i=0;i<points.size();i++){auto p=points[i];out["corners"].push_back({p.x,p.y});centre+=cv::Point2d(p.x,p.y);if(i%cols+1<cols)spacings.push_back(cv::norm(p-points[i+1]));if(i+cols<points.size())spacings.push_back(cv::norm(p-points[i+cols]));}
 auto bounds=cv::boundingRect(points);auto spacing_stats=stats(spacings);
 double minimum=*std::min_element(spacings.begin(),spacings.end());
 bool clipped=bounds.x<3||bounds.y<3||bounds.x+bounds.width>gray.cols-3||bounds.y+bounds.height>gray.rows-3;
 out["area_ratio"]=double(bounds.area())/gray.total();out["minimum_square_spacing_px"]=minimum;out["square_spacing_px"]=spacing_stats;
 out["centre_normalized"]={centre.x/points.size()/gray.cols,centre.y/points.size()/gray.rows};
 cv::Mat lap;cv::Laplacian(gray(bounds),lap,CV_64F);cv::Scalar mean,sd;cv::meanStdDev(lap,mean,sd);out["sharpness_laplacian_variance"]=sd[0]*sd[0];
 out["accepted"]=!clipped&&minimum>=min_spacing;out["reason"]=clipped?"board_clipped":minimum<min_spacing?"corners_too_small_use_larger_board_or_move_closer":"ok";
 return out;
}
json inspect(const fs::path& path,int cols,int rows,double min_spacing){return inspect_image(cv::imread(path.string(),cv::IMREAD_GRAYSCALE),cols,rows,min_spacing);}

void project(const std::vector<cv::Point3f>& obj,const cv::Mat& r,const cv::Mat& t,const cv::Mat& K,const cv::Mat& D,bool fish,std::vector<cv::Point2f>& out){if(fish)cv::fisheye::projectPoints(obj,out,r,t,K,D);else cv::projectPoints(obj,r,t,K,D,out);}
json fit(const std::vector<View>& views,const std::vector<cv::Point3f>& obj,cv::Size size,const std::string& model){
 bool fish=model=="fisheye4";std::vector<std::vector<cv::Point3f>> object_sets;std::vector<std::vector<cv::Point2f>> image_sets;
 for(const auto& v:views)if(v.split=="fit"){object_sets.push_back(obj);image_sets.push_back(v.corners);}
 json result={{"model",model},{"fit_views",image_sets.size()},{"success",false},{"deployment","EXPERIMENTAL ONLY: parameters are nested to prevent loading this as mast intrinsics"}};
 if(image_sets.size()<8){result["error"]="Need at least 8 fit views";return result;}
 cv::Mat K=cv::Mat::eye(3,3,CV_64F),D;std::vector<cv::Mat> rr,tt;
 try{
  double rms;
  auto historical=read("/tmp/elp-extended-calibration-work/baseline-intrinsics.json");
  for(int y=0;y<3;y++)for(int x=0;x<3;x++)K.at<double>(y,x)=historical["camera_matrix"][y][x].get<double>();
  if(fish){D=(cv::Mat_<double>(4,1)<<1./3.,2./15.,17./315.,62./2835.);rms=cv::fisheye::calibrate(object_sets,image_sets,size,K,D,rr,tt,cv::fisheye::CALIB_USE_INTRINSIC_GUESS|cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC|cv::fisheye::CALIB_CHECK_COND|cv::fisheye::CALIB_FIX_SKEW,cv::TermCriteria(3,500,1e-10));}
  else {
   D=cv::Mat::zeros(1,model=="rational8"?historical["dist_coeffs"].size():5,CV_64F);
   if(model=="rational8")for(int x=0;x<D.cols;x++)D.at<double>(0,x)=historical["dist_coeffs"][x].get<double>();
   rms=cv::calibrateCamera(object_sets,image_sets,size,K,D,rr,tt,(model=="rational8"?cv::CALIB_RATIONAL_MODEL:0)|cv::CALIB_USE_LU|cv::CALIB_USE_INTRINSIC_GUESS,cv::TermCriteria(3,500,1e-10));
  }
  result["initialization"]="Independent historical intrinsics K; standard D=0, rational historical D, fisheye tan-series D; no current dataset fitted intrinsics reused across folds";
  if(!cv::checkRange(K)||!cv::checkRange(D)||K.at<double>(0,0)<=0||K.at<double>(1,1)<=0||!std::isfinite(rms))throw std::runtime_error("Nonfinite/invalid fitted parameters");
  result["success"]=true;result["fit_rms_px"]=rms;result["parameters"]={{"K",matrix(K)},{"D",matrix(D.reshape(1,1))}};
  result["active_distortion_coefficients"]=fish?4:model=="rational8"?8:5;
  result["validation_views"]=json::array();std::vector<double> held_errors;
  int attempted=0,failed=0;json bins=json::object();
  for(const auto& v:views)if(v.split=="validation"){
   attempted++;json row={{"id",v.id},{"zone",v.zone},{"depth_band",v.depth},{"success",false}};
   try{
    // Estimate this held-out view's pose from 2/3 of its corners; score the other 1/3.
    std::vector<cv::Point3f> pose_obj;std::vector<cv::Point2f> pose_img;
    for(size_t i=0;i<obj.size();i++)if(i%3!=0){pose_obj.push_back(obj[i]);pose_img.push_back(v.corners[i]);}
    cv::Mat r,t;bool ok;
    if(fish){std::vector<cv::Point2f> normalized;cv::fisheye::undistortPoints(pose_img,normalized,K,D);ok=cv::solvePnP(pose_obj,normalized,cv::Mat::eye(3,3,CV_64F),cv::noArray(),r,t,false,cv::SOLVEPNP_ITERATIVE);}
    else ok=cv::solvePnP(pose_obj,pose_img,K,D,r,t,false,cv::SOLVEPNP_ITERATIVE);
    if(!ok||!cv::checkRange(r)||!cv::checkRange(t))throw std::runtime_error("Held-out board pose failed");
    cv::Mat rotation;cv::Rodrigues(r,rotation);
    for(auto p:obj)if(rotation.at<double>(2,0)*p.x+rotation.at<double>(2,1)*p.y+t.at<double>(2)<=0)throw std::runtime_error("Held-out board is behind camera");
    std::vector<cv::Point2f> pred;project(obj,r,t,K,D,fish,pred);std::vector<double> errors;
    for(size_t i=0;i<obj.size();i++)if(i%3==0){double e=cv::norm(pred[i]-v.corners[i]);if(!std::isfinite(e))throw std::runtime_error("Nonfinite held-out projection");errors.push_back(e);}
    row["success"]=true;row["scored_corners"]=errors.size();row["error_px"]=stats(errors);
    held_errors.insert(held_errors.end(),errors.begin(),errors.end());
   }catch(const std::exception& e){row["error"]=e.what();failed++;}
   result["validation_views"].push_back(row);
  }
  result["validation_attempts"]=attempted;result["validation_failures"]=failed;result["validation_scored_corner_error_px"]=stats(held_errors);
  result["validation_method"]="Intrinsics fitted on fit views only; each validation pose fitted on corners i%3!=0, errors scored on i%3==0 in ORIGINAL image pixels. No failure/outlier silently removed.";
 }catch(const std::exception& e){result["success"]=false;result["error"]=e.what();}
 return result;
}
int run_fit(const fs::path& input,const fs::path& output){
 if(fs::exists(output))throw std::runtime_error("Choose a NEW output folder");auto data=read(input);auto protocol=data["protocol"];
 auto obj=board(protocol["cols"],protocol["rows"],protocol["square_size_mm"]);std::vector<View> views;
 for(auto& value:data["views"]){View v;v.id=value["id"];v.split=value["split"];v.zone=value["zone"];v.depth=value["depth_band"];for(auto& p:value["corners"])v.corners.emplace_back(p[0],p[1]);if(v.corners.size()!=obj.size())throw std::runtime_error("Wrong corner count");views.push_back(v);}
 cv::Size size(data["image_size"][0],data["image_size"][1]);fs::create_directories(output);
 json results={{"format","mast.calibration-study/1"},{"opencv_version",CV_VERSION},{"image_size",data["image_size"]},{"protocol",protocol},{"models",json::array()},{"warning","No production calibration replaced. Fisheye coefficients are NOT compatible with the current mast standard solvePnP/projectPoints path."}};
 for(std::string model:{"pinhole5","rational8","fisheye4"}){auto result=fit(views,obj,size,model);write(output/(model+".json"),result);results["models"].push_back(result);std::cout<<model<<": "<<(result.value("success",false)?"fit completed":"FAILED")<<" | validation "<<result.value("validation_scored_corner_error_px",json(nullptr)).dump()<<std::endl;}
 write(output/"comparison.json",results);return 0;
}
int self_test(){
 auto obj=board(6,9,25.8);cv::Size size(1920,1200);cv::Mat K=(cv::Mat_<double>(3,3)<<650.,0.,965.,0.,660.,598.,0.,0.,1.);
 for(bool fish:{false,true}){
  cv::Mat D=fish?(cv::Mat_<double>(4,1)<<-.05,.003,0.,0.):(cv::Mat_<double>(5,1)<<.08,-.015,.001,-.001,.002);
  std::vector<View> views;
  for(int i=0;i<35;i++){
   double z=600+(i%4)*300.;cv::Mat r=(cv::Mat_<double>(3,1)<<.12*(i%5-2),.15*((i/5)%5-2),.06*(i%3-1));
   cv::Mat t=(cv::Mat_<double>(3,1)<<((i%5)-2)*z*.18-60.,((i/5)%3-1)*z*.2-95.,z);
   View v;v.id=std::to_string(i);v.split=i%5==0?"validation":"fit";v.zone="synthetic";v.depth="synthetic";project(obj,r,t,K,D,fish,v.corners);views.push_back(v);
  }
  auto result=fit(views,obj,size,fish?"fisheye4":"pinhole5");
  if(!result.value("success",false)||result.value("validation_failures",1)!=0||result["validation_scored_corner_error_px"]["rms"].get<double>()>.01)throw std::runtime_error("Synthetic calibration/held-out scoring failed: "+result.dump());
  if(std::abs(result["parameters"]["K"][0][0].get<double>()-650)>1.)throw std::runtime_error("Synthetic focal recovery failed");
  if(!fish){auto rational=fit(views,obj,size,"rational8");if(!rational.value("success",false)||rational.value("validation_failures",1)!=0||rational["validation_scored_corner_error_px"]["rms"].get<double>()>.01)throw std::runtime_error("Synthetic rational validation failed");}
 }
 cv::Mat target(12*40,9*40,CV_8U,cv::Scalar(255));
 for(int y=0;y<10;y++)for(int x=0;x<7;x++)if((x+y)%2==0)cv::rectangle(target,cv::Rect((x+1)*40,(y+1)*40,40,40),cv::Scalar(0),cv::FILLED);
 auto quality=inspect_image(target,6,9,8);
 if(!quality.value("accepted",false)||quality["corners"].size()!=54||std::abs(quality["minimum_square_spacing_px"].get<double>()-40)>1)throw std::runtime_error("Synthetic SB checkerboard test failed");
 if(inspect_image(target,6,9,45).value("accepted",true))throw std::runtime_error("Square-spacing guard failed");
 std::cout<<"PASS three-model fit, focal recovery, withheld-corner scoring, SB detection and square-spacing guard; OpenCV "<<CV_VERSION<<'\n';return 0;
}
int main(int argc,char** argv){try{cv::setNumThreads(1);if(argc==2&&std::string(argv[1])=="--self-test")return self_test();if(argc==7&&std::string(argv[1])=="inspect"){write(argv[3],inspect(argv[2],std::stoi(argv[4]),std::stoi(argv[5]),std::stod(argv[6])));return 0;}if(argc==4&&std::string(argv[1])=="fit")return run_fit(argv[2],argv[3]);std::cerr<<"Usage: calibration-study inspect IMAGE NEW_JSON COLS ROWS MIN_SPACING | fit STUDY_JSON NEW_OUTPUT | --self-test\n";return 2;}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
