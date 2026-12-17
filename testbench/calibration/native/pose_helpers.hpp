#pragma once
// Offline diagnostic: never opens a camera, listener or network connection.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "matvision/aruco.hpp"
#include "matvision/table.hpp"
using nlohmann::json;
namespace fs=std::filesystem;
using Clock=std::chrono::steady_clock;
json read_json(const fs::path& p){std::ifstream f(p); if(!f)throw std::runtime_error("Cannot read "+p.string());json j;f>>j;return j;}
double milliseconds(Clock::time_point a){return std::chrono::duration<double,std::milli>(Clock::now()-a).count();}
struct Pose{cv::Mat r,t;bool ok=false;double ms=0;std::string error;};
std::vector<cv::Point3d> square(double size){double h=size/2;return {{-h,h,0},{h,h,0},{h,-h,0},{-h,-h,0}};}
json describe(const Pose& p,const matvision::Marker& image,double size,double inward,const matvision::Intrinsics& intr,const matvision::TableLocalization& table){
 json j={{"success",p.ok},{"solve_ms",p.ms}};
 if(!p.error.empty())j["error"]=p.error;
 if(!p.ok)return j;
 try{
  if(!cv::checkRange(p.r)||!cv::checkRange(p.t))throw std::runtime_error("nonfinite pose");
  cv::Mat rvec=p.r.reshape(1,3),tvec=p.t.reshape(1,3),r;cv::Rodrigues(rvec,r);
  cv::Vec3d t(tvec.at<double>(0),tvec.at<double>(1),tvec.at<double>(2));
  cv::Mat rotation=table.rotation_t*r;
  cv::Vec3d n(rotation.at<double>(0,2),rotation.at<double>(1,2),rotation.at<double>(2,2));
  auto pos=table.tag_position(rvec,tvec);
  auto centre=table.camera_to_table(t)-n*inward;
  auto object_points=square(size);
  std::vector<cv::Point2d> projected;cv::projectPoints(object_points,rvec,tvec,intr.camera_matrix,intr.dist_coeffs,projected);
  double sum=0;bool positive=true;
  for(size_t i=0;i<image.size();i++){
   double dx=projected[i].x-image[i].x,dy=projected[i].y-image[i].y;sum+=dx*dx+dy*dy;
   const auto& q=object_points[i];
   if(r.at<double>(2,0)*q.x+r.at<double>(2,1)*q.y+t[2]<=0)positive=false;
  }
  double rms=std::sqrt(sum/image.size());
  if(!std::isfinite(rms)||!std::isfinite(pos.x)||!std::isfinite(pos.y)||!std::isfinite(pos.z))throw std::runtime_error("nonfinite result");
  j["marker"]=pos.to_json(8);j["block_center"]={{"x",centre[0]},{"y",centre[1]},{"z",centre[2]}};
  j["rotation_marker_to_table"]=json::array();for(int row=0;row<3;row++)j["rotation_marker_to_table"].push_back({rotation.at<double>(row,0),rotation.at<double>(row,1),rotation.at<double>(row,2)});
  j["normal"]={n[0],n[1],n[2]};j["reprojection_rms_px"]=rms;j["positive_corner_depths"]=positive;
  j["rvec"]={rvec.at<double>(0),rvec.at<double>(1),rvec.at<double>(2)};j["tvec"]={t[0],t[1],t[2]};
 }catch(const std::exception& e){j["success"]=false;j["error"]=e.what();}
 return j;
}
